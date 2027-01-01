# ADS-B receiver: the PC streams 1090 MHz baseband samples (8-bit I/Q at 2.4 Msps, the rtl_sdr
# format) over Ethernet; the board, with no CPU, finds the Mode S replies, checks and corrects
# their CRC, decodes identity, altitude, velocity and position (CPR), keeps a table of 64
# aircraft and draws a live map with flight labels on VGA (Nexys A7). Receive only.
# Guide: docs/learn/91-adsb-receiver.md.
#
#   make model        the model's own checks: CRC and syndromes vs long division, known messages
#                     and CPR pairs, the preamble rule, chunked == whole stream, datagrams (~20 s)
#   make gen          rewrite rtl/ab_tables.svh from model/gen.py (gen-check: compare)
#   make test         the core (magnitude .. tracker .. VGA pins) vs the model bit for bit:
#                     clean, weak, slow feed, overlaps, dense fruit, other settings, busy airspace,
#                     table full, map change; positions at the poles / date line / zone edges,
#                     the 40-bit sample count wrapping (5.3 days); the tracker alone: slot reuse,
#                     the scrub, the 24-bit table time wrapping (7.95 h) (~3 min)
#   make board        the whole board top with a PC on its Ethernet pins, junk datagrams too (~50 s)
#   make formal       the network side (formal/ab_udp): k-induction + covers
#   make eval         decode rate vs SNR and overlaps, false messages, airspace, against
#                     dump1090-fa if built -> model/results.md, results.png (AB_QUICK=1: shorter)
#   make demo         made-up airspace through the model (make demo BOARD=ip: through the board)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv
CORE = $(addprefix rtl/,$(shell cat rtl/adsb.f))

.PHONY: model gen gen-check test board formal eval demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py test_edges.py test_trk.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal ab_udp

eval:
	cd model && $(PY) evaluate.py

demo:
	$(PY) host/ab_host.py demo --seconds 10 $(if $(BOARD),--board $(BOARD),--model)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED -Wno-UNUSEDSIGNAL $(NET) -Irtl -I../chesshw/rtl $(CORE) \
	    rtl/ab_udp.sv board/nexys_a7_ab_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_ab_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash adsb/scripts/est.sh
