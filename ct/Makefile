# Hardware CT scanner: the PC simulates a parallel-beam X-ray scanner (phantoms, photon noise,
# detector gains) and sends each view's photon counts over Ethernet; the board turns counts into line
# integrals, filters two views at a time with the ramp filter on FFTs, backprojects 16 pixels a clock
# into a 256x256 image and shows the picture on VGA as it builds up, all in RTL with no CPU
# (Nexys A7). Guide: docs/learn/85-ct-scanner.md.
#
#   make model        the model's log2, filter, backprojection, display and datagrams vs float
#                     and scikit-image references (~20 s)
#   make gen          rewrite rtl/ct_tables.svh from model/gen.py (make gen-check: compare only)
#   make test         the core vs the model bit for bit: whole scans, pairing rules, settings and
#                     presets, saturation, back-to-back scans, the VGA pins (~40 s)
#   make board        the whole board top with a PC on its Ethernet pins (~30 s)
#   make formal       the display gain divider and the pair buffer control (formal/ct_div, ct_in)
#   make eval         image quality: board vs float vs scikit-image, dose, filters, views,
#                     calibration, metal (~25 s) -> model/results.md, results.png
#   make demo         a head scan through the model (make demo BOARD=ip: the board)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check test board formal eval demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal ct_div ct_in

eval:
	cd model && $(PY) evaluate.py

demo:
	mkdir -p build
	$(PY) host/ct_host.py $(if $(BOARD),demo --board $(BOARD),scan --model --out build/head.png)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl -I../radar/rtl -I../chesshw/rtl $$(sed 's#^#rtl/#' rtl/ct.f) \
	    ../radar/rtl/rd_fft.sv rtl/ct_udp.sv board/nexys_a7_ct_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_ct_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash ct/scripts/est.sh
