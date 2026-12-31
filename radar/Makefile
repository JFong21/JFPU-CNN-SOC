# FMCW radar signal processor: the PC sends the raw ADC samples of a simulated 77 GHz FMCW radar
# (512 samples x 128 chirps a frame) over Ethernet; the board does the range FFT, the corner turn,
# the Doppler FFT, a two-pass log CFAR detector, shows the range-Doppler map with the targets
# marked and listed on VGA, and sends the detections back, all in RTL with no CPU (Nexys A7).
# Guide: docs/learn/84-radar-processor.md.
#
#   make model        the model's FFT vs numpy, the log2, the map vs the float reference, the CFAR,
#                     gen tables, datagrams, the screen text (~1 s)
#   make gen          rewrite rtl/rd_tables.svh from model/gen.py (make gen-check: compare only)
#   make units        the streaming FFT alone vs the model: sizes, scaling, gaps, full scale (~10 s)
#   make test         the core (range, corner turn, Doppler, CFAR, text, VGA) vs the model bit for
#                     bit: whole frames, settings, many targets and clipping, the VGA pins (~30 s)
#   make board        the whole board top with a PC on its Ethernet pins (~20 s)
#   make formal       the FFT stages vs a textbook butterfly + the RAM delay line (formal/rd_fft),
#                     the top-12 list (formal/rd_rank) (~1 min)
#   make eval         false alarms and detection probability vs SNR: the board next to float
#                     detectors, and the street scene (~2 min) -> model/results.md, results.png
#   make demo         the moving street scene through the model (make demo BOARD=ip: the board)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check units test board formal eval demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

units:
	cd dv && $(PY) -m pytest -q test_fft.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal rd_fft rd_rank

eval:
	cd model && $(PY) evaluate.py

demo:
	$(PY) host/rd_host.py demo $(if $(BOARD),--board $(BOARD),--model --frames 20)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl -I../chesshw/rtl $$(sed 's#^#rtl/#' rtl/radar.f) rtl/rd_udp.sv \
	    board/nexys_a7_rd_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_rd_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash radar/scripts/est.sh
